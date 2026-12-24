//! Von Mises plasticity on the Green–Lagrange strain, with its history in
//! the data of each integration point (ChFieldData).
//!
//! The multiphysics framework ships no plastic stress material. This one
//! uses only the hooks the framework defines for it:
//! CreateMaterialPointData gives each point its plastic strain εp,
//! ComputeStress runs the return map of ChContinuumPlasticVonMises on the
//! elastic guess E − εp and keeps the result as a trial, and
//! ComputeUpdateEndStep commits the trial. The tangent is the derivative of
//! the return map, so yielding does not slow a Newton loop; [VonMisesPlastic::with_elastic_tangent] keeps the elastic C that a
//! class derived from ChMaterial3DStressStVenant inherits.
//!
//! The point data hold εp in engineering Voigt order xx, yy, zz, xy, yz,
//! xz (the order of `plasticity`), so shear entries are twice the tensor
//! components.

use super::{Elastic, Error, Matrix3, Modulus, Voigt};
use crate::plasticity::{State, VonMises};

/// Values per point of one plastic material: εp in engineering order.
pub const PLASTIC_WIDTH: usize = 6;

/// Largest flow, relative to the elastic guess, that the tangent takes for
/// rounding of a point on the yield surface.
const FLOW_ROUNDING: f64 = 1e-10;

/// St Venant–Kirchhoff elasticity with von Mises flow on E − εp and no
/// hardening.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct VonMisesPlastic {
    elastic: Elastic,
    yield_strain: f64,
    elastic_tangent: bool,
}

impl VonMisesPlastic {
    /// The elastic constants and a positive equivalent yield strain; the
    /// yield stress is 2 μ times this strain, as in
    /// ChContinuumPlasticVonMises.
    pub fn new(elastic: Elastic, yield_strain: f64) -> Result<Self, Error> {
        let m = Self {
            elastic,
            yield_strain,
            elastic_tangent: false,
        };
        m.law()?;
        Ok(m)
    }

    /// Use the elastic C as the tangent whatever the history, the
    /// ComputeTangentModulus that ChMaterial3DStressStVenant hands down to a
    /// plastic class: Newton loops then take several times as many solves while
    /// points yield.
    pub fn with_elastic_tangent(mut self, on: bool) -> Self {
        self.elastic_tangent = on;
        self
    }

    /// Whether [Self::with_elastic_tangent] is on.
    pub fn elastic_tangent(&self) -> bool {
        self.elastic_tangent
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

    /// The return map of the elastic guess E − εp at the right Cauchy–Green
    /// tensor C and the committed plastic strain εp.
    fn return_map(
        &self,
        c: &Matrix3,
        committed: &[f64],
    ) -> Result<(State, [f64; PLASTIC_WIDTH]), Error> {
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
        Ok((state, *committed))
    }

    /// ComputeStress from the right Cauchy–Green tensor C and the committed
    /// plastic strain; returns S and the trial plastic strain.
    pub(super) fn stress(
        &self,
        c: &Matrix3,
        committed: &[f64],
    ) -> Result<(Voigt, [f64; 6]), Error> {
        let (state, committed) = self.return_map(c, committed)?;
        let s = state.stress;
        let trial = std::array::from_fn(|i| committed[i] + state.plastic[i]);
        if !trial.iter().all(|v: &f64| v.is_finite()) {
            return Err(Error::InvalidDeformation);
        }
        Ok((ORDER.map(|i| s[i]), trial))
    }

    /// ComputeTangentModulus: dS / dE of the return map at a fixed history,
    /// `K 1⊗1 + 2 μ θ P_dev − 2 μ θ n⊗n` with `θ = R / |s_trial|` where the
    /// point yields (`plasticity::State::tangent`) and the elastic C elsewhere.
    /// A point that committed its flow lies on the yield surface to rounding;
    /// a flow below [FLOW_ROUNDING] of the elastic guess counts as none, so
    /// that rounding does not choose the branch.
    pub(super) fn tangent(&self, c: &Matrix3, committed: &[f64]) -> Result<Modulus, Error> {
        if self.elastic_tangent {
            return Ok(self.elastic.stress_strain_matrix());
        }
        let (state, _) = self.return_map(c, committed)?;
        let largest = |v: [f64; 6]| v.iter().fold(0f64, |m, x| m.max(x.abs()));
        if largest(state.plastic) <= FLOW_ROUNDING * largest(state.strain) {
            return Ok(self.elastic.stress_strain_matrix());
        }
        Ok(ORDER.map(|i| ORDER.map(|j| state.tangent[i][j])))
    }
}

/// The places of the field Voigt order xx, yy, zz, yz, xz, xy in the order
/// xx, yy, zz, xy, yz, xz of `plasticity`.
const ORDER: [usize; 6] = [0, 1, 2, 4, 5, 3];
