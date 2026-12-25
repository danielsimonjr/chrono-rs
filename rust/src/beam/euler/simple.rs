//! `ChBeamSectionEulerSimple` and `ChBeamSectionRayleighSimple`: a uniform section by its area and moments.
use super::{positive, GenericSection, Placement, Section, Shape};
use crate::beam::SectionMass;

/// A centered section of one material. The rigidities are E A, G J, E Iyy and E Izz.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SimpleSection {
    /// `SetArea` in m².
    pub area: f64,
    /// `SetIyy` in m⁴, for flexion about Y.
    pub iyy: f64,
    /// `SetIzz` in m⁴, for flexion about Z.
    pub izz: f64,
    /// `SetJ`: the torsion constant in m⁴.
    pub j: f64,
    /// `SetKsy`: the Timoshenko shear factor along Y. The Euler beam does not use the shear factors.
    pub ksy: f64,
    /// `SetKsz`: the Timoshenko shear factor along Z.
    pub ksz: f64,
    /// Young modulus in Pa.
    pub young: f64,
    /// Shear modulus in Pa.
    pub shear: f64,
    /// Density in kg/m³.
    pub density: f64,
    /// Mass-proportional Rayleigh damping in 1/s.
    pub alpha: f64,
    /// Stiffness-proportional Rayleigh damping in s.
    pub beta: f64,
    /// `SetArtificialJyyJzzFactor` in m²; see [`SectionMass::artificial_inertia`].
    pub artificial_inertia: f64,
    /// `ChBeamSectionRayleighSimple`: rotary inertia about Y and Z and gyroscopic torque.
    pub rayleigh: bool,
}

impl Default for SimpleSection {
    /// The C++ defaults: a square of 10 mm, E = 10 MPa, Poisson ratio 0.3, 1000 kg/m³ and the stiffness damping 0.01.
    fn default() -> Self {
        let mut section = Self {
            area: 0.,
            iyy: 0.,
            izz: 0.,
            j: 0.,
            ksy: 0.,
            ksz: 0.,
            young: 1e7,
            shear: 1e7 / 2.6,
            density: 1000.,
            alpha: 0.,
            beta: 0.01,
            artificial_inertia: SectionMass::ARTIFICIAL_INERTIA,
            rayleigh: false,
        };
        let shape = Shape::Rectangular {
            width_y: 0.01,
            width_z: 0.01,
        };
        section.set_shape(shape).expect("square section");
        section
    }
}

impl SimpleSection {
    /// `SetAsRectangularSection` and `SetAsCircularSection`: the area, the moments and the shear factors of Timoshenko and
    /// Gere for the present Poisson ratio E / 2G - 1. Refused, unchanged, for a size or a modulus that is not positive.
    pub fn set_shape(&mut self, shape: Shape) -> Option<()> {
        let (area, iyy, izz, j) = shape.moments()?;
        let poisson = self.young / (2. * self.shear) - 1.;
        let ks = match shape {
            Shape::Rectangular { .. } => 10. * (1. + poisson) / (12. + 11. * poisson),
            Shape::Circular { .. } => 6. * (1. + poisson) / (7. + 6. * poisson),
        };
        if ![self.young, self.shear].into_iter().all(positive) || !ks.is_finite() {
            return None;
        }
        *self = Self {
            area,
            iyy,
            izz,
            j,
            ksy: ks,
            ksz: ks,
            ..*self
        };
        Some(())
    }

    /// `SetShearModulusFromPoisson`: G = E / (2 (1 + ν)). The shear factors stay. Refused, unchanged, unless ν > -1.
    pub fn set_shear_from_poisson(&mut self, poisson: f64) -> Option<()> {
        let shear = self.young / (2. * (1. + poisson));
        positive(shear).then(|| self.shear = shear)
    }

    /// Whether an element accepts the section: positive finite values, and damping and artificial inertia not negative.
    pub fn is_valid(&self) -> bool {
        self.generic(Placement::default()).is_some()
    }

    /// The rigidities and the mass of the section for [`super::MemberSection::Generic`], with the placement of
    /// `ChBeamSectionEulerAdvanced`. `None` for invalid values.
    pub fn generic(&self, placement: Placement) -> Option<GenericSection> {
        let Self { area, density, .. } = *self;
        let sizes = [area, self.iyy, self.izz, self.j, self.ksy, self.ksz];
        let laws = [self.young, self.shear, density];
        let loose = [self.alpha, self.beta, self.artificial_inertia];
        if !sizes.into_iter().chain(laws).all(positive)
            || !loose.into_iter().all(|x| x.is_finite() && x >= 0.)
        {
            return None;
        }
        let (jyy, jzz) = (self.iyy * density, self.izz * density);
        let section = GenericSection {
            ea: area * self.young,
            gj: self.j * self.shear,
            eiy: self.iyy * self.young,
            eiz: self.izz * self.young,
            mass: SectionMass {
                mass_per_length: area * density,
                polar_inertia_per_length: jyy + jzz,
                mass_center: [0.; 2],
                transverse_inertia_per_length: self.rayleigh.then_some([jyy, jzz, 0.]),
                artificial_inertia: self.artificial_inertia,
                quadratic_terms: self.rayleigh,
            },
            placement,
            alpha: self.alpha,
            beta: self.beta,
        };
        let mass = section.mass;
        [section.ea, section.gj, section.eiy, section.eiz]
            .into_iter()
            .chain([mass.mass_per_length, mass.polar_inertia_per_length])
            .all(positive)
            .then_some(section)
    }

    /// The section of a shape with the moduli, the density and the damping of `section`; `None` for invalid ones.
    pub fn uniform(section: Section) -> Option<Self> {
        let mut simple = Self {
            young: section.young,
            shear: section.shear,
            density: section.density,
            alpha: section.alpha,
            beta: section.beta,
            ..Self::default()
        };
        simple.set_shape(section.shape)?;
        Some(simple)
    }
}
