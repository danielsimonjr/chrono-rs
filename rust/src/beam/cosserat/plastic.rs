// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! Local return mapping for ChPlasticityCosseratLumped with linear hardening.
use super::{apply, Matrix, Section};

/// Constants for the six cut resultants, ordered axial, shear Y/Z,
/// torsion, bending Y/Z. Isotropic hardening increases each yield limit
/// with accumulated flow. Kinematic hardening shifts the yield surface
/// with signed plastic strain. All three arrays are nonnegative.
///
/// Chrono's Y shear branch tests for negative excess before iterating
/// while excess is positive, so this component stays elastic even above
/// its limit. This model reproduces that behavior. The remaining channels
/// are processed once in order, with no coupled yield surface.
#[derive(Clone, Copy, Debug)]
pub struct Plasticity {
    pub yield_limits: [f64; 6],
    pub isotropic: [f64; 6],
    pub kinematic: [f64; 6],
    pub tolerance: f64,
    pub max_iterations: usize,
}

impl Default for Plasticity {
    fn default() -> Self {
        Self {
            yield_limits: [1000.; 6],
            isotropic: [0.; 6],
            kinematic: [0.; 6],
            tolerance: 1e-7,
            max_iterations: 5,
        }
    }
}

/// History of a single material point. Start unloaded with Default.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PlasticState {
    accumulated: [f64; 6],
    plastic: [f64; 6],
}

impl PlasticState {
    /// Signed plastic strains and curvatures.
    pub fn plastic(self) -> [f64; 6] {
        self.plastic
    }

    /// Accumulated flow `p_strain_acc` of `ChBeamMaterialInternalData`:
    /// the sum of the six accumulators, entry 0 of the checkpoint.
    pub fn accumulated_flow(self) -> f64 {
        self.accumulated.into_iter().sum()
    }

    /// Accumulated absolute increments per component.
    pub fn accumulated(self) -> [f64; 6] {
        self.accumulated
    }

    /// The thirteen numeric entries of ChInternalDataLumpedCosserat:
    /// total accumulated flow, six accumulators, six signed strains.
    pub fn checkpoint(self) -> [f64; 13] {
        let mut block = [0.; 13];
        block[0] = self.accumulated_flow();
        block[1..7].copy_from_slice(&self.accumulated);
        block[7..].copy_from_slice(&self.plastic);
        block
    }

    pub fn from_checkpoint(block: [f64; 13]) -> Option<Self> {
        let state = Self {
            accumulated: block[1..7].try_into().ok()?,
            plastic: block[7..].try_into().ok()?,
        };
        (state.valid() && block[0] == state.accumulated.into_iter().sum::<f64>()).then_some(state)
    }

    fn valid(self) -> bool {
        self.accumulated.into_iter().sum::<f64>().is_finite()
            && self
                .accumulated
                .into_iter()
                .zip(self.plastic)
                .all(|(a, p)| p.abs() <= a)
    }
}

/// Candidate stress and history. Damping is a separate contribution.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PlasticTrial {
    /// Local cut force followed by local cut torque.
    pub stress: [f64; 6],
    pub elastic: [f64; 6],
    pub state: PlasticState,
}

impl Plasticity {
    pub fn is_valid(self) -> bool {
        (1..=1000).contains(&self.max_iterations)
            && self
                .yield_limits
                .into_iter()
                .chain(self.isotropic)
                .chain(self.kinematic)
                .chain([self.tolerance])
                .all(|x| x.is_finite() && x >= 0.)
    }

    /// Compute a return from a frozen incoming history without changing it.
    /// Like Chrono, use the secant stress/elastic strain in each channel
    /// and update all stresses after each correction. Singular corrections,
    /// non-finite results and exhaustion of the iteration budget fail.
    pub fn trial(
        &self,
        section: &Section,
        mut state: PlasticState,
        strain: [f64; 6],
    ) -> Option<PlasticTrial> {
        if !self.is_valid() {
            return None;
        }
        let mut elastic = std::array::from_fn(|i| strain[i] - state.plastic[i]);
        let mut stress = apply(section.stiffness(), elastic)?;
        // The original Y-shear guard cannot enter the positive excess loop.
        for i in [0, 2, 3, 4, 5] {
            let mut gamma = 0.;
            let mut iterations = 0;
            loop {
                let limit = self.yield_limits[i] + self.isotropic[i] * state.accumulated[i];
                let eta = stress[i] - self.kinematic[i] * state.plastic[i];
                let excess = eta.abs() - limit;
                if !excess.is_finite() {
                    return None;
                }
                if excess <= self.tolerance {
                    break;
                }
                if iterations == self.max_iterations {
                    return None;
                }
                let tangent = stress[i] / elastic[i] + (self.kinematic[i] + self.isotropic[i]);
                if !tangent.is_finite() || tangent <= 0. || stress[i] == 0. {
                    return None;
                }
                let previous = gamma;
                gamma += excess / tangent;
                let increment = gamma - previous;
                let signed = increment.copysign(stress[i]);
                state.accumulated[i] += increment;
                state.plastic[i] += signed;
                elastic[i] -= signed;
                stress = apply(section.stiffness(), elastic)?;
                iterations += 1;
            }
        }
        state.valid().then_some(PlasticTrial {
            stress,
            elastic,
            state,
        })
    }

    /// Commit a successful trial. Failure leaves the point unchanged.
    pub fn advance(
        &self,
        section: &Section,
        state: &mut PlasticState,
        strain: [f64; 6],
    ) -> Option<PlasticTrial> {
        let trial = self.trial(section, *state, strain)?;
        *state = trial.state;
        Some(trial)
    }

    /// `ChPlasticityCosserat::ComputeStiffnessMatrixElastoplastic`: the
    /// forward-difference elastoplastic stiffness about a trial, with a
    /// strain step of 1e-6. All seven evaluations start from the same
    /// incoming history. When the trial needs no return mapping, the
    /// elastic matrix of `section`, as the C++ documentation states. With
    /// `compiled_quirks` the forward differences run below yield too, as
    /// in compiled Chrono, whose lumped return mapping reports a return
    /// always (ChBeamSectionCosserat.cpp:800).
    pub fn stiffness(
        &self,
        section: &Section,
        state: PlasticState,
        mut strain: [f64; 6],
        compiled_quirks: bool,
    ) -> Option<Matrix> {
        let trial = self.trial(section, state, strain)?;
        if !compiled_quirks && trial.state == state {
            return Some(*section.stiffness());
        }
        let base = trial.stress;
        let mut k = [[0.; 6]; 6];
        for i in 0..6 {
            strain[i] += 1e-6;
            let next = self.trial(section, state, strain)?.stress;
            for j in 0..6 {
                k[j][i] = (next[j] - base[j]) * 1e6;
            }
            strain[i] -= 1e-6;
        }
        k.as_flattened().iter().all(|x| x.is_finite()).then_some(k)
    }
}
