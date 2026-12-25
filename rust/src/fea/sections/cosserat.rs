// Copyright (c) 2014 projectchrono.org. BSD license, see LICENSE.
//! `ChBeamSectionCosserat`: one elastic law with its damping, an inertia
//! and an optional plasticity, as used by `ChElementBeamIGA`.

use super::{BeamSection, SectionShape};
use crate::beam::{
    cosserat::{Axes, Damping, Inertia, Matrix, PlasticState, Plasticity, Section},
    euler::Shape,
};

/// `ChBeamSectionCosserat`. The damping is part of the elastic
/// [`Section`]; a missing plasticity keeps the section elastic.
#[derive(Clone, Debug)]
pub struct CosseratSection {
    base: BeamSection,
    elasticity: Section,
    inertia: Inertia,
    plasticity: Option<Plasticity>,
}

impl CosseratSection {
    /// `ChBeamSectionCosserat(inertia, elasticity, plasticity)`. Rejects a
    /// plasticity whose limits or iteration budget are invalid.
    pub fn new(
        inertia: Inertia,
        elasticity: Section,
        plasticity: Option<Plasticity>,
    ) -> Option<Self> {
        if plasticity.is_some_and(|p| !p.is_valid()) {
            return None;
        }
        Some(Self {
            base: BeamSection::default(),
            elasticity,
            inertia,
            plasticity,
        })
    }

    fn easy(
        shape: Shape,
        young: f64,
        shear: f64,
        density: f64,
        draw: SectionShape,
    ) -> Option<Self> {
        let elasticity = Section::solid(shape, young, shear, Axes::default(), Damping::default())?;
        let mut section = Self::new(Inertia::solid(shape, density)?, elasticity, None)?;
        section.base.set_draw_shape(draw);
        Some(section)
    }

    /// `ChBeamSectionCosseratEasyRectangular(width_y, width_z, E, G, density)`:
    /// widths in m, moduli in Pa, density in kg/m³.
    pub fn easy_rectangular(
        width_y: f64,
        width_z: f64,
        young: f64,
        shear: f64,
        density: f64,
    ) -> Option<Self> {
        let draw = SectionShape::rectangular(width_y, width_z)?;
        Self::easy(
            Shape::Rectangular { width_y, width_z },
            young,
            shear,
            density,
            draw,
        )
    }

    /// `ChBeamSectionCosseratEasyCircular(diameter, E, G, density)`, drawn
    /// as a circle of ten segments.
    pub fn easy_circular(diameter: f64, young: f64, shear: f64, density: f64) -> Option<Self> {
        let draw = SectionShape::circular(diameter / 2., SectionShape::DEFAULT_RESOLUTION)?;
        Self::easy(Shape::Circular { diameter }, young, shear, density, draw)
    }

    /// The `ChBeamSection` part with the drawing profile.
    pub fn base(&self) -> &BeamSection {
        &self.base
    }
    pub fn base_mut(&mut self) -> &mut BeamSection {
        &mut self.base
    }
    /// `GetElasticity` (and `GetDamping` through [`Section::damping_law`]).
    pub fn elasticity(&self) -> &Section {
        &self.elasticity
    }
    /// `SetElasticity`, also `SetDamping`: the damping belongs to the law.
    pub fn set_elasticity(&mut self, elasticity: Section) {
        self.elasticity = elasticity;
    }
    /// `GetInertia`.
    pub fn inertia(&self) -> Inertia {
        self.inertia
    }
    /// `SetInertia`.
    pub fn set_inertia(&mut self, inertia: Inertia) {
        self.inertia = inertia;
    }
    /// `GetPlasticity`.
    pub fn plasticity(&self) -> Option<Plasticity> {
        self.plasticity
    }
    /// `SetPlasticity`; `None` removes it. An invalid law leaves the section
    /// unchanged and returns `None`.
    pub fn set_plasticity(&mut self, plasticity: Option<Plasticity>) -> Option<()> {
        if plasticity.is_some_and(|p| !p.is_valid()) {
            return None;
        }
        self.plasticity = plasticity;
        Some(())
    }

    /// `ComputeStress`: the elastic cut force and torque, or the return
    /// mapping from `state` when the section has a plasticity and a state
    /// is given. Returns the stress and the updated history.
    pub fn stress(
        &self,
        strain: [f64; 6],
        state: Option<PlasticState>,
    ) -> Option<([f64; 6], Option<PlasticState>)> {
        match (self.plasticity, state) {
            (Some(law), Some(state)) => {
                let t = law.trial(&self.elasticity, state, strain)?;
                Some((t.stress, Some(t.state)))
            }
            _ => {
                let r = self.elasticity.evaluate(strain, [0.; 6])?;
                Some((
                    [
                        r.force.x, r.force.y, r.force.z, r.torque.x, r.torque.y, r.torque.z,
                    ],
                    state,
                ))
            }
        }
    }

    /// `ComputeStiffnessMatrix`: the elastic tangent, or the elastoplastic
    /// one about `state`. Below yield the elastoplastic tangent is the
    /// elastic one, as documented; `compiled_quirks` gives the forward
    /// differences of compiled Chrono there (see [`Plasticity::stiffness`]).
    pub fn stiffness(
        &self,
        strain: [f64; 6],
        state: Option<PlasticState>,
        compiled_quirks: bool,
    ) -> Option<Matrix> {
        match (self.plasticity, state) {
            (Some(law), Some(state)) => {
                law.stiffness(&self.elasticity, state, strain, compiled_quirks)
            }
            _ => Some(*self.elasticity.stiffness()),
        }
    }
}
